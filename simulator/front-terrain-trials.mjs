// Reproduce the paired compact FS90 terrain trials with the shipped ESP32 controller.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import crypto from 'node:crypto';
import {fileURLToPath} from 'node:url';
import {execFileSync} from 'node:child_process';
import init from '@mujoco/mujoco';
import {Run,RAD,HOME} from './src/physics.mjs';
import {profiles,smoothTable} from './src/school-drives.mjs';
import {createTerrainController} from './src/terrain-control.mjs';
const mj=await init();
const round=(v,d=3)=>Number(v.toFixed(d));
const hash=p=>crypto.createHash('sha256').update(fs.readFileSync(new URL(p,import.meta.url))).digest('hex');
const legs=['front_left','front_right','rear_left','rear_right'];
const ids=['smooth','front','cruise','high','adaptive'];
const frac=(xs,p)=>[...xs].sort((a,b)=>a-b)[Math.floor((xs.length-1)*p)];
function caseSpec(course,level,seed=42,friction=.65,offset=0,sensor='exact'){
  return {course,level,seed,friction,approach_offset_mm:offset,sensor};
}
function noise(seed){
  return ()=>{seed=(1664525*seed+1013904223)>>>0;return 2*(seed/4294967296)-1;};
}
function trial(spec,id='adaptive',seconds=20,trace=null,command=()=>[1,0]){
  const random=noise(spec.seed+47012);
  const custom=['cruise','high','adaptive'].includes(id);
  const policy=custom?createTerrainController({ablation:id}):null;
  const observed=custom?{
    reset(){policy.reset();},
    tick(sample){
      let hips=Array.from(sample.hips);
      if(spec.sensor==='noisy')hips=hips.map(v=>Math.round(v+random()));
      if(spec.sensor==='offset')hips=hips.map((v,i)=>Math.round((v+(i?-.8:.8))*2)/2);
      const out=policy.tick({...sample,hips});
      if(trace)trace.push({hips,d:sample.direction,t:sample.turn,q:[...out],state:policy.state,cycles:policy.cycles,switches:policy.switches});
      return out;
    }
  }:null;
  const drive=id==='smooth'?{...profiles.front,gaitTable:smoothTable}:profiles.front;
  const r=new Run(mj,spec.course,spec.level,spec.friction,spec.seed,drive,id==='front'?'feedback':false,true,observed);
  const m=r.model,d=r.data;
  try {
    if(spec.approach_offset_mm){const dx=spec.approach_offset_mm/1000;d.qpos[0]+=dx;r.startX+=dx;mj.mj_forward(m,d);}
    const pad=legs.map((_,i)=>mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM.value,'pad'+i));
    assert.ok(pad.every(id=>id>=0));
    const peak=[0,0,0,0],positions=legs.map(()=>[]),excursions=legs.map(()=>[]);
    const liftCycle=legs.map(()=>({onGround:false,swingPeak:0,offSince:null}));
    let finish=null,highTicks=0,maxSide=0,highSince=null,maxSlew=0;
    let old=HOME;
    const entries=[];
    for(let k=0;k<seconds*500 && !r.fallen;k++){
      const [dn,turn]=command(k*.002);
      r.tick(id==='front'?1.15:.95,dn,turn);
      if(policy?.state){highTicks++;if(highSince===null){highSince=r.time;entries.push(round(r.time));}}else highSince=null;
      if(k%10===0){
        const targets=Array.from(d.ctrl,x=>x/RAD);
        maxSlew=Math.max(maxSlew,...targets.map((v,i)=>Math.abs(v-old[i])));
        old=targets;maxSide=Math.max(maxSide,Math.abs(d.qpos[1]));
      }
      if(k%10===9 && finish===null && legs.every((_,i)=>d.site_xpos[3*i]>.4 && Math.abs(d.site_xpos[3*i+1])<.30))finish=r.time;
      if(spec.course==='flat' && r.time>=1 && r.time<=8){
        for(let i=0;i<4;i++){
          const g=pad[i];
          // Exact lower support point of the tilted spherical-ended pad against flat z=0.
          const mm=1000*(d.geom_xpos[3*g+2]-m.geom_size[3*g]-Math.abs(d.geom_xmat[9*g+8])*m.geom_size[3*g+1]);
          const foot=liftCycle[i],loaded=d.sensordata[i]>.03;
          peak[i]=Math.max(peak[i],mm);
          if(!loaded){
            positions[i].push(mm);
            if(foot.onGround){foot.offSince=r.time;foot.swingPeak=0;}
            foot.swingPeak=Math.max(foot.swingPeak,mm);
          }else if(!foot.onGround && foot.offSince!==null){
            if(r.time-foot.offSince>.06)excursions[i].push(foot.swingPeak);
            foot.offSince=null;
          }
          foot.onGround=loaded;
        }
      }
    }
    if(custom)assert.ok(maxSlew<7.00001,'Command slew exceeded');
    const limited=r.joints.map(j=>100*j.limited/r.ticks);
    const row={x_mm:round(1000*(d.qpos[0]-r.startX),1),all_feet_up_s:r.crossedAt===null?null:round(r.crossedAt),
      finish_s:r.finishAt??null,corridor_400mm_s:finish,fell:r.fallen,yaw_deg:round(r.yawTravel,1),peak_tilt_deg:round(r.worstTilt,1),
      peak_nm:round(r.peakTorque,6),rms_max_nm:round(Math.max(...r.joints.map(j=>Math.sqrt(j.squares/r.ticks))),6),
      max_limited_pct:round(Math.max(...limited),1),limited_pct:limited.map(n=>round(n,1)),max_slew_deg_20ms:round(maxSlew,2),
      switches:policy?.switches??null,high_s:policy?round(highTicks*.002,2):null,
      first_high_s:entries[0]??null,maximum_side_mm:round(maxSide*1000,1)};
    if(spec.course==='flat')row.sole_height_mm={peak:peak.map(x=>round(x,1)),swing_p95:positions.map(xs=>round(frac(xs,.95)??0,1)),
      median_stride_peak:excursions.map(xs=>xs.length?round(frac(xs,.5),1):null),complete_swings:excursions.map(xs=>xs.length)};
    return row;
  }finally{r.dispose();}
}
function passed(spec,r){
  if(r.fell)return false;
  if(spec.course==='step')return r.all_feet_up_s!==null;
  if(spec.course==='home')return r.all_feet_up_s!==null&&r.finish_s!==null;
  return r.corridor_400mm_s!==null;
}
// Geometry seeds affect yard and rocks only. Steps and ramps use independent
// starting distances and friction values to create genuinely different physical trials.
const nominal=[caseSpec('flat',0),caseSpec('home',15),caseSpec('yard',5),caseSpec('step',18),
  ...[4,8,12,15,20,22].map(h=>caseSpec('step',h)),caseSpec('ramp',8),caseSpec('rocks',8)];
const withheld=[];
for(const [seed,mu,off] of [[137,.57,-7],[263,.69,5],[401,.74,-3],[587,.61,8],[811,.67,-5],[1109,.72,2]]){
  for(const [course,h] of [['step',12],['step',15],['step',18],['home',15],['yard',7],['rocks',10],['ramp',9]])
    withheld.push(caseSpec(course,h,seed,mu,off));
}
function matrix(specs){return specs.map(s=>({conditions:s,results:Object.fromEntries(ids.map(id=>[id,trial(s,id)]))}));}
function summaries(rows){
  return Object.fromEntries(['all','step','home','yard','rocks','ramp'].map(course=>{
    const set=rows.filter(r=>course==='all'||r.conditions.course===course);
    return [course,{n:set.length,...Object.fromEntries(ids.map(id=>[id,set.filter(r=>passed(r.conditions,r.results[id])).length]))}];
  }));
}
const canonicalRows=matrix(nominal);
const canonical=Object.fromEntries(canonicalRows.slice(0,4).map(r=>[r.conditions.course,r.results.adaptive]));
const held=matrix(withheld);
const sensor=nominal.slice(0,4).flatMap(spec=>['exact','noisy','offset'].map(kind=>{
  const s={...spec,sensor:kind};return {conditions:s,result:trial(s)};
}));
const trace=[];
trial(caseSpec('step',18),'adaptive',20,trace);
trial(caseSpec('flat',0),'adaptive',8,trace,s=>s<2?[1,1]:s<4?[0,-1]:s<6?[-1,0]:[0,0]);
function parity(){
  const dir=fs.mkdtempSync(path.join(os.tmpdir(),'compact-terrain-parity-'));
  try{
    const cpp=path.join(dir,'check.cpp'),exe=path.join(dir,'check');
    fs.writeFileSync(cpp,`#include "TerrainGait.h"
#include <cstdio>
int main(){
  TerrainGait p; int index=0,d,t;float left,right;
  while(std::scanf("%d%d%f%f",&d,&t,&left,&right)==4) {
    if(index==0||index==1000)p.reset(); ++index; p.tick(left,right,d,t);
    std::printf("%d %d %d",p.state(),p.cycles(),p.switches());
    for(int j=0;j<8;++j) std::printf(" %.4f",p.target(j));
    std::puts("");
  }
}`);
    execFileSync(process.env.CXX??'c++',['-O2','-std=c++17','-I',fileURLToPath(new URL('../firmware/RoboDogTest/',import.meta.url)),cpp,'-o',exe]);
    const input=trace.map(x=>[x.d,x.t,...x.hips].join(' ')).join('\n');
    const lines=execFileSync(exe,[],{input,encoding:'utf8'}).trim().split('\n');
    assert.equal(lines.length,trace.length);
    let worst=0;
    lines.forEach((s,i)=>{
      const [state,cycles,switches,...q]=s.split(' ').map(Number),sample=trace[i];
      assert.deepEqual([state,cycles,switches],[sample.state,sample.cycles,sample.switches]);
      q.forEach((v,j)=>{worst=Math.max(worst,Math.abs(v-sample.q[j]));});
    });
    assert.ok(worst<.00001);
    return {native_vs_wasm_frames:lines.length,joints:8,max_command_error_deg:round(worst,9),states_cycles_entries_matched:true,
      sources:['20 s measured hips approaching the 18 mm step','8 s measured turn, pivot, reverse, stop with second independent reset']};
  }finally{fs.rmSync(dir,{recursive:true,force:true});}
}
const report={
 schema:1,model:'MuJoCo 4.0.1 simulation; physical robot unbuilt',mass_g:profiles.front.mass,supply_v:5,
 channels:legs.flatMap(l=>[l+'_hip',l+'_knee']),solve_dt_s:.002,controller_dt_s:.02,horizon_s:20,links_mm:[40,35],
 stall_nm:profiles.front.stall,working_cap_nm:profiles.front.cap,no_load_seconds_per_60deg:profiles.front.seconds60,
 algorithms:{smooth:'Legacy smooth joint table, 0.95 Hz; 196 g controlled comparison',front:'Previous two-hip feedback gait at its original 1.15 Hz; identical 196 g physics',cruise:'New cruise fixed, detector disabled',high:'New recovery trajectory fixed from start',adaptive:'Shipped binary: phase-conditioned two-hip residual, switched trajectories'},
 metrics:{inputs:'Only two front measured hip angles, operator direction/turn and the 20 ms clock are passed to the new gait.',
   pass:'step requires all feet inside plateau and each loaded >=0.03 N within preceding 1.5 s. Home additionally requires all feet past x=400 mm in +/-300 mm corridor; other terrain requires that same 400 mm gate without a fall by 20 s.',
   finish_s:'The UI finish is defined for home/yard. corridor_400mm_s measures the same gate for every route.',
   clearance:'True bottom of each oriented capsule on flat floor, sampled 500 Hz between 1 and 8 s. Entries in leg order. Median stride peak uses complete swings exceeding 60 ms.',
   load:'Moments at the MuJoCo actuator. limited_pct counts time when requested PD effort exceeds speed-dependent directional bound, including braking. These are not motor currents.',
   observation:'noisy uses deterministic independent uniform [-1,+1] degree per hip plus rounding to 1 degree. offset uses +0.8/-0.8 deg per hip and quantization to 0.5 degrees.',
   selection:'Cruise phase and excursion, recovery path, phase-dependent nominal errors and detector were selected in simulation. Search used geometry seeds 17, 42, 83 and variations of approach to known steps. Six withheld seeds and their paired friction/start offsets were excluded from tuning.'},
 controller_sha256:Object.fromEntries(['../firmware/RoboDogTest/TerrainGait.h','../firmware/RoboDogTest/TerrainGaitTables.h','./src/terrain-policy-bytes.mjs','./src/terrain-gait-design.json','./src/physics.mjs'].map(p=>[p,hash(p)])),
 parity:parity(),canonical,nominal:canonicalRows,heldout_summary:summaries(held),heldout:held,sensor_trials:sensor,
 maneuvers:Object.fromEntries([['left_pivot',0,1],['right_pivot',0,-1],['left_arc',1,1],['right_arc',1,-1],['back',-1,0]].map(([name,d,t])=>[name,trial(caseSpec('flat',0),'adaptive',8,null,()=>[d,t])]))};
assert.ok(report.canonical.step.all_feet_up_s!==null);
assert.equal(report.canonical.flat.switches,0);
assert.ok(report.maneuvers.left_pivot.yaw_deg>30 && report.maneuvers.right_pivot.yaw_deg< -30);
fs.writeFileSync(new URL('../checks/front_terrain.json',import.meta.url),JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({canonical,heldout:report.heldout_summary,parity:report.parity},null,2));
